# Set one encoder's zero: the joint's current position becomes its URDF
# zero, kept in the board's flash. Host -> firmware, topic ~/zero_joint,
# RELIABLE. Contract version 2.
#
# BARC sends it only after asking "are you sure?" and an explicit yes, from
# the Status tab, beside the encoder's angle (EncoderState). The firmware
# obeys it only with the arm disarmed (not every driver ordered on: J2 and
# J3 may still hold it after a stop, or drivers be on by hand) and the CAN
# bus up; what it did is reported in EncoderState.zero_seq and
# zero_result. The node's own buttons do the same by hand: ONE button held
# 2 s, disarmed and with the CAN bus up (two at once set nothing; E1+E6 is
# the tool's safe mode).
# J4's encoder is on the motor: its zero also resets the motor turn count
# kept in flash.

uint8 joint               # 1..6
uint32 seq                # grows with every order; the same seq again is
                          # the same order, a lower one is ignored
