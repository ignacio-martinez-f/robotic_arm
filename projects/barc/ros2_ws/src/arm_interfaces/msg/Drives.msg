# The host's order to turn the arm's drives on or off: the power-on protocol.
# Host -> firmware, topic ~/drives of the firmware's node, RELIABLE.
#
# NOT YET IN THE FIRMWARE (2026-11-27): defined here, with arm_control's side
# (its ~/set_drives service), for the firmware to implement. Until it does,
# arm_control answers that the arm does not take the order, and the arm cannot
# be enabled from BARC over USB or WiFi. Adding it means rebuilding the
# firmware's micro-ROS library with this package (test_contract.py). The
# firmware's plan (projects/barc/firmware/PLAN.md, Stage 3) makes it per
# driver, for the Status tab's Advanced section.
#
# The firmware boots with its drives OFF: an arm that comes up powered would
# hold, or jump to, whatever its first sample says. They go on only when the
# host asks (on: true), and off when it asks (on: false), when the host's
# Estop engages, when the button is pressed, and when the host goes silent
# for 3 s or the CAN bus to the encoders' node does (the emergency stop:
# braked first, then every drive but J2 and J3 cut).
# After a stop is released they stay OFF until asked again: the arm may have
# moved under its own weight, and the host sends it HOME after enabling.
#
# Not an ExecCommand and not the Estop: a STOP is about a trajectory and the
# Estop about an emergency, while this is the arm's ordinary on and off. Off
# from here is not urgent and goes with the ramp: the host only sends it with
# the arm at rest in its rest posture.
#
# WHICH DRIVES is the firmware's policy, as for the Estop; never in this
# message.
#
# REPEATED like the Estop: while on, the host sends it again twice a second, so
# a firmware that rebooted or reconnected does not stay powered by an order it
# no longer has, nor unpowered by one it lost. What the arm does about it is
# reported in ExecStatus.energised.

bool on                   # true: drives on. false: drives off.

uint32 seq                # grows with every new order, also across restarts
                          # of the host's node; an order with a lower seq
                          # than the last one obeyed is ignored, as for the
                          # Estop. The same seq again is the same order.
