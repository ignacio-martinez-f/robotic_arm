# What the ARM says is wrong with itself. Firmware -> host, topic /arm_fault,
# RELIABLE, on change. With the simulator, system_watchdog publishes it when
# a fault is injected (~/simulate_arm_fault).
#
# Contract version 2: moved here from barc_interfaces, so that this package
# is the whole contract between the arm and BARC, and with fixed sizes (no
# std_msgs/Header, no strings): micro-ROS allocates statically. The joint
# is a number; the words are the host's.
#
# It names the fault. It does not carry the measurement behind it, and that
# is the point: the thresholds are FIRMWARE POLICY, for the same reason the
# list of joints to de-energise is. The firmware holds the sensor and has to
# act on it whether or not ROS is listening.
#
# So system_watchdog does not compute any of this. It receives the fault and
# turns it into the alarm the rest of the system understands -- the same
# shape as /estop_button, where the arm reports and ROS reflects.
#
# Published ON CHANGE, and FAULT_NONE clears. Silence is not "no fault": it
# is nobody having said anything, which is what a missing link looks like.

uint8 FAULT_NONE=0
uint8 FAULT_TILT_WARN=1       # off level enough to spoil the work    -> HALT
uint8 FAULT_TILT_CRITICAL=2   # going over                      -> DEENERGISE
uint8 FAULT_ENCODER_LOST=3    # one joint has no reading              -> HALT
uint8 FAULT_ENCODER_BUS=4     # the node reading them went quiet      -> HALT
uint8 FAULT_DRIVER=5          # a driver that should be on is not     -> HALT
uint8 FAULT_FOLLOWING=6       # a joint does not follow its order: moved,
                              # its encoder does not see it; the firmware has
                              # made a silent stop (ExecStatus.STOP_FOLLOWING)
                              #                                       -> HALT
uint8 fault

uint8 joint                   # which joint, 1..6, when the fault is about
                              # one; 0 otherwise
