# What each encoder reads, before it becomes a joint angle, and what became
# of the last ZeroJoint. Firmware -> host, topic ~/encoders, RELIABLE, 5 Hz
# and when a zero or a mode is set. Contract version 2; the control modes,
# version 3.
#
# For BARC's Status tab: each encoder's angle beside its joint, the joint's
# control mode, and the "set zero" button. /joint_states stays the arm's position (corrected,
# with J4 through its turn count); this is the sensor itself. Encoders are
# on the joint's output for J1, J2, J3, J5 and on the motor for J4 and J6.

float32[6] angle          # rad, each encoder's own angle minus its zero,
                          # in [-pi, pi); joint_1..joint_6
uint8 valid               # bit j (0..5): encoder j+1 is reading; an angle
                          # whose bit is clear means nothing

uint32 zero_seq           # the seq of the last ZeroJoint handled (0: none)
uint8 ZERO_NONE=0         # none handled since boot
uint8 ZERO_DONE=1         # set and saved to flash
uint8 ZERO_REFUSED_ARMED=2    # refused: the arm is moving. BARC decides
                              # when a zero may be set (master-slave, the
                              # owner, 2026-12-01); the board refuses only
                              # what it cannot do
uint8 ZERO_REFUSED_ENCODER=3  # refused: that encoder is not reading
uint8 ZERO_REFUSED_CAN=4      # refused: the CAN bus to the node is down
uint8 ZERO_REFUSED_JOINT=5    # refused: no such joint
uint8 zero_result

# The control mode per joint (contract 3): bit j (0..5) = joint j+1.
uint8 closed_loop         # configured closed loop (ControlMode, the
                          # `closed_loop` key); clear: open loop
uint8 closed_active       # running closed loop now: configured closed, its
                          # encoder reading and its zero saved. A joint
                          # configured closed runs open loop while one of
                          # those is missing; the mock reports the configured

uint32 mode_seq           # the seq of the last ControlMode handled (0: none)
uint8 MODE_NONE=0         # none handled since boot
uint8 MODE_DONE=1         # saved to flash and running
uint8 MODE_REFUSED_ARMED=2    # refused: the arm is moving (a flash write
                              # would hold its steps back)
uint8 MODE_REFUSED_FLASH=3    # refused: the flash could not be written
uint8 mode_result
