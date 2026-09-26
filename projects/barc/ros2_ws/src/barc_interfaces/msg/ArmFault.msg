# What the ARM says is wrong with itself. Published by the arm's firmware over
# USB and WiFi; with the simulator, by system_watchdog when a fault is injected
# (~/simulate_arm_fault).
#
# It names the fault. It does not carry the measurement behind it, and that is
# the point: the thresholds are FIRMWARE POLICY, for the same reason the list of
# joints to de-energise is. The firmware holds the sensor and has to act on it
# whether or not ROS is listening, so a tilt limit living in a ROS parameter
# would be a second opinion that is wrong exactly when it matters.
#
# So system_watchdog does not compute any of this. It receives the fault and
# turns it into the alarm the rest of the system understands -- the same shape
# as /estop_button, where the arm reports and ROS reflects.
#
# Published ON CHANGE, and FAULT_NONE clears. Silence is not "no fault": it is
# nobody having said anything, which is what a missing link looks like.

std_msgs/Header header

uint8 FAULT_NONE=0
uint8 FAULT_TILT_WARN=1       # off level enough to spoil the work    -> HALT
uint8 FAULT_TILT_CRITICAL=2   # going over                      -> DEENERGISE
uint8 FAULT_ENCODER_LOST=3    # one joint has no reading              -> HALT
uint8 FAULT_ENCODER_BUS=4     # the node reading them went quiet      -> HALT
uint8 FAULT_DRIVER=5          # a driver that should be on is not     -> HALT
uint8 fault

string joint      # which joint, when the fault is about one. Empty otherwise.
string detail     # the firmware's own words, if it has any. Optional: the
                  # watchdog writes a usable message either way.
